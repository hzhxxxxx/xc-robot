#!/usr/bin/env python3
"""
简化版手眼标定 - 专门针对纯平移应用优化
核心思路：忽略旋转矩阵，只计算平移偏移量
适用于：机械臂末端只做平移运动，不改变姿态的场景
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

class SimplifiedHandEyeCalibration:
    def __init__(self, board_width=418.0, board_height=340.0):
        """
        初始化简化版手眼标定 - 专为纯平移优化
        
        Args:
            board_width: 标定板宽度 (mm)
            board_height: 标定板高度 (mm)
        """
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
        self.output_dir = os.path.join(current_dir, "biaoding_translation_only")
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
    
    def detect_calibration_board_center(self, image_path: str) -> Tuple[bool, Optional[np.ndarray]]:
        """
        检测标定板中心点
        简化版：只找到标定板中心，不需要所有角点
        
        Returns:
            (是否找到, 中心点坐标)
        """
        image = cv_imread_unicode(image_path)
        if image is None:
            return False, None
            
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        
        # 白色区域提取
        _, white_mask = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY)
        
        # 形态学操作
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_OPEN, kernel)
        white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_CLOSE, kernel)
        
        # 查找轮廓
        contours, _ = cv2.findContours(white_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if not contours:
            return False, None
        
        # 找到最大的轮廓（应该是标定板）
        largest_contour = max(contours, key=cv2.contourArea)
        
        # 计算轮廓的中心点
        M = cv2.moments(largest_contour)
        if M["m00"] == 0:
            return False, None
        
        center_x = int(M["m10"] / M["m00"])
        center_y = int(M["m01"] / M["m00"])
        
        # 可视化
        vis_image = image.copy()
        cv2.drawContours(vis_image, [largest_contour], -1, (0, 255, 0), 2)
        cv2.circle(vis_image, (center_x, center_y), 10, (0, 0, 255), -1)
        
        image_name = os.path.basename(image_path).replace('.png', '')
        vis_path = os.path.join(self.output_dir, f"{image_name}_center_detection.png")
        cv2.imwrite(vis_path, vis_image)
        
        return True, np.array([center_x, center_y], dtype=np.float32)
    
    def calculate_camera_to_board_translation(self, pixel_center: np.ndarray, board_depth_mm: float) -> np.ndarray:
        """
        计算标定板中心在相机坐标系中的3D位置
        简化假设：标定板平行于相机平面
        """
        # 将像素坐标转换为相机坐标系
        fx, fy = self.camera_matrix[0, 0], self.camera_matrix[1, 1]
        cx, cy = self.camera_matrix[0, 2], self.camera_matrix[1, 2]
        
        # 转换为相机坐标系（单位：米）
        z = board_depth_mm / 1000.0
        x = (pixel_center[0] - cx) * z / fx
        y = (pixel_center[1] - cy) * z / fy
        
        return np.array([x, y, z])
    
    def calibrate_translation_only(self, image_folder: str, board_depth_mm: float = 500.0) -> np.ndarray:
        """
        执行简化版手眼标定 - 只计算平移
        
        Args:
            image_folder: 标定图像文件夹
            board_depth_mm: 标定板到相机的距离 (mm)
            
        Returns:
            平移偏移量 [dx, dy, dz] mm
        """
        print(f"开始简化版手眼标定（纯平移）")
        print(f"标定板深度设定为: {board_depth_mm} mm")
        
        # 查找所有标定图像
        image_files = []
        for filename in os.listdir(image_folder):
            if filename.endswith(('.png', '.jpg', '.jpeg')) and '[' in filename:
                image_files.append(filename)
        
        if len(image_files) < 2:
            raise ValueError(f"需要至少2张标定图像，当前只有{len(image_files)}张")
        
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
            ret, center_pixel = self.detect_calibration_board_center(image_path)
            if not ret:
                continue
            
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
                    'translation_offset': translation_offset
                })
                
                print(f"处理成功: {filename}")
                print(f"  相机位置: {camera_pos * 1000} mm")
                print(f"  机械臂位置: {robot_pos * 1000} mm")
                print(f"  平移偏移: {translation_offset * 1000} mm")
                
            except Exception as e:
                print(f"处理失败 {filename}: {e}")
                continue
        
        if len(translation_samples) < 2:
            raise ValueError(f"有效数据不足，需要至少2组，当前只有{len(translation_samples)}组")
        
        # 计算平均平移偏移量
        all_offsets = np.array([sample['translation_offset'] for sample in translation_samples])
        avg_translation = np.mean(all_offsets, axis=0)
        
        # 计算标准差，评估一致性
        std_translation = np.std(all_offsets, axis=0)
        
        print(f"\n🎉 简化版手眼标定完成！")
        print(f"使用{len(translation_samples)}组有效数据")
        print(f"平均平移偏移量 (mm): {avg_translation * 1000}")
        print(f"标准差 (mm): {std_translation * 1000}")
        print(f"一致性评估: {'良好' if np.all(std_translation * 1000 < 50) else '较差，建议重新采集数据'}")
        
        # 保存结果
        self.save_calibration_results(avg_translation, translation_samples)
        
        return avg_translation
    
    def save_calibration_results(self, translation_offset: np.ndarray, samples: List):
        """保存标定结果"""
        # 转换为毫米
        translation_mm = translation_offset * 1000.0
        
        # 保存numpy数组
        np.save(os.path.join(self.output_dir, 'translation_only_calibration.npy'), translation_mm)
        
        # 保存文本结果
        result_path = os.path.join(self.output_dir, 'translation_only_result.txt')
        
        with open(result_path, 'w', encoding='utf-8') as f:
            f.write("简化版手眼标定结果（纯平移）\n")
            f.write("="*60 + "\n\n")
            
            f.write("🎯 标定特点：\n")
            f.write("- 专门针对纯平移应用优化\n")
            f.write("- 忽略旋转关系，只计算平移偏移\n")
            f.write("- 适用于机械臂末端只做平移运动的场景\n\n")
            
            f.write("📐 标定参数：\n")
            f.write(f"- 标定板尺寸: {self.board_width}mm × {self.board_height}mm\n")
            f.write(f"- 标定板深度: 500mm (固定值)\n")
            f.write(f"- 有效数据组数: {len(samples)}\n\n")
            
            f.write("🔧 标定结果：\n")
            f.write(f"平移偏移量 (mm): [{translation_mm[0]:.1f}, {translation_mm[1]:.1f}, {translation_mm[2]:.1f}]\n\n")
            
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
                f.write(f"  相机位置: {sample['camera_pos'] * 1000} mm\n")
                f.write(f"  机械臂位置: {sample['robot_pos'] * 1000} mm\n")
                f.write(f"  平移偏移: {sample['translation_offset'] * 1000} mm\n\n")
            
            f.write(f"标定时间: {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        
        print(f"\n🎉 标定结果已保存到: {result_path}")
        print(f"平移偏移量: {translation_mm} mm")

def main():
    """主函数"""
    # 创建简化版标定器
    calibrator = SimplifiedHandEyeCalibration(
        board_width=418.0,
        board_height=340.0
    )
    
    # 图像文件夹路径
    image_folder = r"C:\Users\Administrator\Desktop\相机图片标定板"
    
    try:
        # 执行简化版标定
        translation_offset = calibrator.calibrate_translation_only(
            image_folder, 
            board_depth_mm=500.0  # 标定板到相机的距离
        )
        
        print(f"\n🎯 简化版手眼标定成功完成！")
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