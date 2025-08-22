#!/usr/bin/env python3
"""
改进版手眼标定 - 修复标定板识别问题
核心改进：优化标定板检测算法，提高识别精度
"""

import cv2
import numpy as np
import os
import re
from typing import List, Tuple, Optional
import shutil
import time

def cv_imread_unicode(filepath):
    """解决OpenCV无法读取包含中文路径的图像问题"""
    try:
        with open(filepath, 'rb') as f:
            data = f.read()
        data = np.frombuffer(data, dtype=np.uint8)
        image = cv2.imdecode(data, cv2.IMREAD_COLOR)
        return image
    except Exception as e:
        print(f"读取图像失败: {filepath}, 错误: {e}")
        return None

class ImprovedHandEyeCalibration:
    def __init__(self, board_width=418.0, board_height=340.0):
        """初始化改进版手眼标定"""
        self.board_width = board_width
        self.board_height = board_height
        
        # 相机内参
        self.camera_matrix = np.array([
            [1027.17, 0, 960],
            [0, 1032.69, 540],
            [0, 0, 1]
        ], dtype=np.float32)
        
        # 畸变参数
        self.dist_coeffs = np.array([
            -0.018, 0.003, 0.0, 0.0, 0.0
        ], dtype=np.float32)
        
        # 输出文件夹
        current_dir = os.path.dirname(os.path.abspath(__file__))
        self.output_dir = os.path.join(current_dir, "biaoding_improved")
        self._setup_output_directory()
    
    def _setup_output_directory(self):
        """设置输出目录"""
        if os.path.exists(self.output_dir):
            shutil.rmtree(self.output_dir)
        os.makedirs(self.output_dir, exist_ok=True)
        print(f"创建输出目录: {self.output_dir}")
    
    def parse_pose_from_filename(self, filename: str) -> Optional[np.ndarray]:
        """从文件名中解析机械臂位姿 [x, y, z, rx, ry, rz]"""
        pattern = r'\[([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+)\]'
        match = re.search(pattern, filename)
        
        if match:
            pose = [float(x) for x in match.groups()]
            return np.array(pose)
        return None
    
    def detect_calibration_board_center_improved(self, image_path: str) -> Tuple[bool, Optional[np.ndarray], Optional[np.ndarray]]:
        """
        改进的标定板中心检测算法
        结合圆形检测和轮廓分析，提高精度
        
        Returns:
            (是否找到, 中心点坐标, 调试图像)
        """
        image = cv_imread_unicode(image_path)
        if image is None:
            return False, None, None
            
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        
        # 方法1：改进的圆形检测
        center_method1 = self._detect_center_with_circles(gray, image.copy())
        
        # 方法2：基于圆形网格检测
        center_method2 = self._detect_center_with_grid(gray, image.copy())
        
        # 选择最佳结果
        centers = []
        if center_method1 is not None:
            centers.append(center_method1)
        if center_method2 is not None:
            centers.append(center_method2)
        
        if not centers:
            # 保存失败图像用于调试
            debug_image = image.copy()
            cv2.putText(debug_image, "Detection Failed", (50, 50), 
                       cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            return False, None, debug_image
        
        # 计算平均中心点
        final_center = np.mean(centers, axis=0)
        
        # 创建可视化图像
        vis_image = image.copy()
        cv2.circle(vis_image, tuple(final_center.astype(int)), 15, (0, 0, 255), -1)
        cv2.circle(vis_image, tuple(final_center.astype(int)), 20, (255, 255, 255), 2)
        
        # 标记检测到的中心点
        for i, center in enumerate(centers):
            color = (0, 255, 0) if i == 0 else (255, 0, 0)
            cv2.circle(vis_image, tuple(center.astype(int)), 10, color, 2)
            cv2.putText(vis_image, f"M{i+1}", tuple(center.astype(int)), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
        
        return True, final_center.astype(np.float32), vis_image
    
    def _detect_center_with_circles(self, gray, debug_image):
        """使用圆形检测算法找中心"""
        # 白色区域提取
        _, white_mask = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY)
        
        # 形态学操作
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_OPEN, kernel)
        white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_CLOSE, kernel)
        
        # 多参数组HoughCircles检测
        param_sets = [
            (1, 30, 50, 25, 10, 35),   # 大圆参数
            (1, 40, 60, 30, 12, 40),   # 更大圆参数
            (1, 25, 40, 20, 8, 30),    # 中等圆参数
            (2, 50, 70, 35, 15, 45),   # dp=2参数
        ]
        
        best_circles = None
        best_count = 0
        
        for dp, minDist, param1, param2, minR, maxR in param_sets:
            circles = cv2.HoughCircles(
                white_mask, cv2.HOUGH_GRADIENT,
                dp=dp, minDist=minDist,
                param1=param1, param2=param2,
                minRadius=minR, maxRadius=maxR
            )
            
            if circles is not None:
                circles = np.round(circles[0, :]).astype("int")
                
                # 过滤白色圆形
                filtered_circles = []
                for (x, y, r) in circles:
                    center_region = gray[max(0, y-r//2):min(gray.shape[0], y+r//2), 
                                        max(0, x-r//2):min(gray.shape[1], x+r//2)]
                    if center_region.size > 0 and center_region.mean() > 180:
                        filtered_circles.append((x, y, r))
                
                if len(filtered_circles) >= 15:  # 至少15个圆
                    if len(filtered_circles) > best_count:
                        best_circles = filtered_circles
                        best_count = len(filtered_circles)
        
        if best_circles is not None and len(best_circles) >= 15:
            # 计算所有检测到的圆形的中心
            all_centers = np.array([(x, y) for x, y, r in best_circles])
            center = np.mean(all_centers, axis=0)
            return center
        
        return None
    
    def _detect_center_with_grid(self, gray, debug_image):
        """使用网格检测算法找中心"""
        # 使用原有的圆形网格检测代码（从hand_eye_calibration_opencv_fixed.py）
        # 白色区域提取
        _, white_mask = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY)
        
        # 形态学操作
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_OPEN, kernel)
        white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_CLOSE, kernel)
        
        # 高斯模糊
        blurred = cv2.GaussianBlur(white_mask, (5, 5), 0)
        
        # HoughCircles检测
        circles = cv2.HoughCircles(
            blurred, cv2.HOUGH_GRADIENT,
            dp=1, minDist=40, param1=60, param2=30,
            minRadius=12, maxRadius=40
        )
        
        if circles is not None:
            circles = np.round(circles[0, :]).astype("int")
            
            # 过滤白色圆形
            filtered_circles = []
            for (x, y, r) in circles:
                center_region = gray[max(0, y-r//2):min(gray.shape[0], y+r//2), 
                                    max(0, x-r//2):min(gray.shape[1], x+r//2)]
                if center_region.size > 0 and center_region.mean() > 180:
                    filtered_circles.append((x, y, r))
            
            if len(filtered_circles) >= 15:
                # 计算所有圆形的中心
                all_centers = np.array([(x, y) for x, y, r in filtered_circles])
                center = np.mean(all_centers, axis=0)
                return center
        
        return None
    
    def calculate_camera_to_board_translation(self, pixel_center: np.ndarray, board_depth_mm: float) -> np.ndarray:
        """计算标定板中心在相机坐标系中的3D位置"""
        # 将像素坐标转换为相机坐标系
        fx, fy = self.camera_matrix[0, 0], self.camera_matrix[1, 1]
        cx, cy = self.camera_matrix[0, 2], self.camera_matrix[1, 2]
        
        # 转换为相机坐标系（单位：米）
        z = board_depth_mm / 1000.0
        x = (pixel_center[0] - cx) * z / fx
        y = (pixel_center[1] - cy) * z / fy
        
        return np.array([x, y, z])
    
    def calibrate_improved(self, image_folder: str, board_depth_mm: float = 500.0) -> np.ndarray:
        """执行改进版手眼标定"""
        print(f"开始改进版手眼标定")
        print(f"标定板深度设定为: {board_depth_mm} mm")
        
        # 查找所有标定图像
        image_files = []
        for filename in os.listdir(image_folder):
            if filename.endswith(('.png', '.jpg', '.jpeg')) and '[' in filename:
                image_files.append(filename)
        
        if len(image_files) < 3:
            raise ValueError(f"需要至少3张标定图像，当前只有{len(image_files)}张")
        
        print(f"找到{len(image_files)}张标定图像")
        
        # 收集所有有效的数据
        translation_samples = []
        
        for filename in image_files:
            image_path = os.path.join(image_folder, filename)
            
            # 解析机械臂位姿
            pose = self.parse_pose_from_filename(filename)
            if pose is None:
                continue
            
            # 检测标定板中心
            ret, center_pixel, debug_image = self.detect_calibration_board_center_improved(image_path)
            if not ret:
                print(f"检测失败: {filename}")
                continue
            
            # 保存调试图像
            image_name = os.path.basename(filename).replace('.png', '')
            debug_path = os.path.join(self.output_dir, f"{image_name}_detection.png")
            cv2.imwrite(debug_path, debug_image)
            
            try:
                # 计算标定板在相机坐标系中的位置
                camera_pos = self.calculate_camera_to_board_translation(center_pixel, board_depth_mm)
                
                # 机械臂末端位置（mm）
                robot_pos = pose[:3] / 1000.0  # 转换为米
                
                # 计算平移偏移量：相机位置 -> 机械臂位置
                translation_offset = robot_pos - camera_pos
                
                translation_samples.append({
                    'filename': filename,
                    'camera_pos': camera_pos,
                    'robot_pos': robot_pos,
                    'translation_offset': translation_offset,
                    'center_pixel': center_pixel
                })
                
                print(f"处理成功: {filename}")
                print(f"  检测中心: {center_pixel}")
                print(f"  相机位置: {camera_pos * 1000} mm")
                print(f"  机械臂位置: {robot_pos * 1000} mm")
                print(f"  平移偏移: {translation_offset * 1000} mm")
                
            except Exception as e:
                print(f"处理失败 {filename}: {e}")
                continue
        
        if len(translation_samples) < 3:
            raise ValueError(f"有效数据不足，需要至少3组，当前只有{len(translation_samples)}组")
        
        # 数据一致性检查
        all_offsets = np.array([sample['translation_offset'] for sample in translation_samples])
        
        # 计算统计信息
        mean_translation = np.mean(all_offsets, axis=0)
        std_translation = np.std(all_offsets, axis=0)
        
        # 移除异常值（超过2个标准差的）
        valid_indices = []
        for i, offset in enumerate(all_offsets):
            if np.all(np.abs(offset - mean_translation) <= 2 * std_translation):
                valid_indices.append(i)
        
        if len(valid_indices) < len(translation_samples):
            print(f"移除异常值: {len(translation_samples) - len(valid_indices)} 个")
            translation_samples = [translation_samples[i] for i in valid_indices]
            all_offsets = np.array([sample['translation_offset'] for sample in translation_samples])
            mean_translation = np.mean(all_offsets, axis=0)
            std_translation = np.std(all_offsets, axis=0)
        
        print(f"\n🎉 改进版手眼标定完成！")
        print(f"使用{len(translation_samples)}组有效数据")
        print(f"平均平移偏移量 (mm): {mean_translation * 1000}")
        print(f"标准差 (mm): {std_translation * 1000}")
        print(f"一致性评估: {'优秀' if np.all(std_translation * 1000 < 20) else '良好' if np.all(std_translation * 1000 < 50) else '较差'}")
        
        # 保存结果
        self.save_calibration_results(mean_translation, translation_samples, std_translation)
        
        return mean_translation
    
    def save_calibration_results(self, translation_offset: np.ndarray, samples: List, std_translation: np.ndarray):
        """保存标定结果"""
        # 转换为毫米
        translation_mm = translation_offset * 1000.0
        std_mm = std_translation * 1000.0
        
        # 保存numpy数组
        np.save(os.path.join(self.output_dir, 'improved_calibration.npy'), translation_mm)
        
        # 保存文本结果
        result_path = os.path.join(self.output_dir, 'improved_result.txt')
        
        with open(result_path, 'w', encoding='utf-8') as f:
            f.write("改进版手眼标定结果\n")
            f.write("="*60 + "\n\n")
            
            f.write("🎯 标定特点：\n")
            f.write("- 改进的标定板检测算法\n")
            f.write("- 多方法融合提高检测精度\n")
            f.write("- 异常值过滤提高结果稳定性\n\n")
            
            f.write("📐 标定参数：\n")
            f.write(f"- 标定板尺寸: {self.board_width}mm × {self.board_height}mm\n")
            f.write(f"- 标定板深度: 500mm (固定值)\n")
            f.write(f"- 有效数据组数: {len(samples)}\n\n")
            
            f.write("🔧 标定结果：\n")
            f.write(f"平移偏移量 (mm): [{translation_mm[0]:.1f}, {translation_mm[1]:.1f}, {translation_mm[2]:.1f}]\n")
            f.write(f"标准差 (mm): [{std_mm[0]:.1f}, {std_mm[1]:.1f}, {std_mm[2]:.1f}]\n\n")
            
            f.write("💡 使用方法：\n")
            f.write("1. 检测到物体在相机坐标系中的位置 (mm)\n")
            f.write("2. 加上此平移偏移量，得到机械臂末端位置\n")
            f.write("3. 机械臂移动到该位置，保持姿态不变\n\n")
            
            f.write("Python代码示例：\n")
            f.write("```python\n")
            f.write("import numpy as np\n\n")
            f.write("# 加载标定结果\n")
            f.write("translation_offset = np.array([")
            f.write(f"{translation_mm[0]:.1f}, {translation_mm[1]:.1f}, {translation_mm[2]:.1f}")
            f.write("])  # mm\n\n")
            f.write("# 使用示例\n")
            f.write("camera_position = np.array([x_cam, y_cam, z_cam])  # mm\n")
            f.write("robot_position = camera_position + translation_offset\n")
            f.write("```\n\n")
            
            f.write("📊 详细数据：\n")
            for i, sample in enumerate(samples):
                f.write(f"样本{i+1} ({sample['filename']}):\n")
                f.write(f"  检测中心: {sample['center_pixel']}\n")
                f.write(f"  相机位置: {sample['camera_pos'] * 1000} mm\n")
                f.write(f"  机械臂位置: {sample['robot_pos'] * 1000} mm\n")
                f.write(f"  平移偏移: {sample['translation_offset'] * 1000} mm\n\n")
            
            f.write(f"标定时间: {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        
        print(f"\n🎉 标定结果已保存到: {result_path}")
        print(f"平移偏移量: {translation_mm} mm")
        print(f"标准差: {std_mm} mm")

def main():
    """主函数"""
    # 创建改进版标定器
    calibrator = ImprovedHandEyeCalibration(
        board_width=418.0,
        board_height=340.0
    )
    
    # 图像文件夹路径
    image_folder = r"C:\Users\Administrator\Desktop\相机图片标定板"
    
    try:
        # 执行改进版标定
        translation_offset = calibrator.calibrate_improved(
            image_folder, 
            board_depth_mm=500.0  # 标定板到相机的距离
        )
        
        print(f"\n🎯 改进版手眼标定成功完成！")
        print(f"💡 使用方法：")
        print(f"   1. 检测物体在相机中的位置 (mm)")
        print(f"   2. 加上平移偏移量: {translation_offset * 1000} mm")
        print(f"   3. 机械臂移动到该位置（保持姿态不变）")
        
    except Exception as e:
        print(f"标定失败: {e}")
        import traceback
        traceback.print_exc()

if __name__ == "__main__":
    main()