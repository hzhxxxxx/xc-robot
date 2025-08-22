#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
使用现有标定照片进行EasyHandEye标定
直接处理用户提供的标定图像，从文件名中提取机械臂位姿
"""

import cv2
import numpy as np
import os
import re
from typing import List, Tuple, Optional
import json
from datetime import datetime
from easy_hand_eye_calibration import EasyHandEyeCalibrator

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

class ExistingImagesCalibrator:
    """使用现有标定照片进行EasyHandEye标定"""
    
    def __init__(self, calibration_mode='AX=ZB'):
        """
        初始化标定器
        
        Args:
            calibration_mode: 标定模式 'AX=XB' 或 'AX=ZB'
        """
        self.calibrator = EasyHandEyeCalibrator(calibration_mode=calibration_mode)
        self.calibration_mode = calibration_mode
        
        print(f"🚀 现有图像EasyHandEye标定器初始化完成")
        print(f"📊 标定模式: {calibration_mode}")
    
    def parse_pose_from_filename(self, filename: str) -> Optional[np.ndarray]:
        """
        从文件名中解析机械臂位姿
        
        Args:
            filename: 文件名，格式如 "[186.4, -11.9, -466.8, 93.7, 49.5, -70.2]_Color.png"
            
        Returns:
            位姿数组 [x, y, z, rx, ry, rz] 或 None
        """
        # 支持多种格式的位姿提取
        patterns = [
            r'\[([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+)\]',
            r'\[([-+]?\d*\.?\d+)\s+([-+]?\d*\.?\d+)\s+([-+]?\d*\.?\d+)\s+([-+]?\d*\.?\d+)\s+([-+]?\d*\.?\d+)\s+([-+]?\d*\.?\d+)\]'
        ]
        
        for pattern in patterns:
            match = re.search(pattern, filename)
            if match:
                pose = [float(x) for x in match.groups()]
                return np.array(pose)
        
        return None
    
    def find_calibration_images(self, image_folder: str) -> List[str]:
        """
        查找标定图像
        
        Args:
            image_folder: 图像文件夹路径
            
        Returns:
            找到的标定图像路径列表
        """
        if not os.path.exists(image_folder):
            raise ValueError(f"图像文件夹不存在: {image_folder}")
        
        image_files = []
        all_files = os.listdir(image_folder)
        
        for filename in all_files:
            if filename.lower().endswith(('.png', '.jpg', '.jpeg', '.bmp')):
                # 检查文件名中是否包含位姿信息
                if '[' in filename and ']' in filename:
                    full_path = os.path.join(image_folder, filename)
                    if os.path.exists(full_path):
                        # 尝试解析位姿
                        pose = self.parse_pose_from_filename(filename)
                        if pose is not None:
                            image_files.append(full_path)
                            print(f"✓ 找到标定图像: {filename}")
                            print(f"  位姿: {pose}")
                        else:
                            print(f"⚠️ 无法解析位姿: {filename}")
        
        return image_files
    
    def calibrate_with_existing_images(self, image_folder: str) -> bool:
        """
        使用现有标定图像进行标定
        
        Args:
            image_folder: 图像文件夹路径
            
        Returns:
            是否标定成功
        """
        print(f"🔍 搜索标定图像...")
        image_files = self.find_calibration_images(image_folder)
        
        if len(image_files) < 3:
            print(f"❌ 标定图像不足: 需要至少3张，找到{len(image_files)}张")
            return False
        
        print(f"📊 找到 {len(image_files)} 张标定图像")
        
        # 处理每张图像
        success_count = 0
        for i, image_path in enumerate(image_files):
            print(f"\n{'='*60}")
            print(f"📸 处理图像 {i+1}/{len(image_files)}")
            print(f"📁 文件: {os.path.basename(image_path)}")
            print(f"{'='*60}")
            
            # 从文件名中提取位姿
            filename = os.path.basename(image_path)
            pose = self.parse_pose_from_filename(filename)
            
            if pose is None:
                print(f"❌ 无法从文件名解析位姿: {filename}")
                continue
            
            # 将位姿转换为字符串格式
            pose_str = f"[{pose[0]:.1f}, {pose[1]:.1f}, {pose[2]:.1f}, {pose[3]:.1f}, {pose[4]:.1f}, {pose[5]:.1f}]"
            
            # 添加标定数据对
            if self.calibrator.add_calibration_pair(image_path, pose_str):
                success_count += 1
                print(f"✅ 标定数据对添加成功 ({success_count}/{len(image_files)})")
            else:
                print(f"❌ 标定数据对添加失败")
        
        print(f"\n📊 数据收集完成:")
        print(f"   成功处理: {success_count} 张图像")
        print(f"   失败处理: {len(image_files) - success_count} 张图像")
        
        if success_count < 3:
            print(f"❌ 有效标定数据不足: {success_count}/3")
            return False
        
        # 执行标定
        print(f"\n🔧 开始{self.calibration_mode}手眼标定...")
        if self.calibrator.calibrate():
            print(f"✅ 标定成功!")
            
            # 显示标定结果
            print(f"\n📊 标定结果:")
            print(f"变换矩阵:")
            print(self.calibrator.hand_eye_transform)
            
            # 验证标定结果
            validation = self.calibrator.validate_calibration()
            print(f"\n📊 验证结果:")
            for key, value in validation.items():
                if key != 'error':
                    print(f"   {key}: {value}")
            
            return True
        else:
            print(f"❌ 标定失败")
            return False
    
    def save_calibration_report(self, output_path: str = None):
        """保存标定报告"""
        if output_path is None:
            output_path = os.path.join(self.calibrator.output_dir, "calibration_report.md")
        
        report = f"""# EasyHandEye标定报告

## 标定信息
- **标定模式**: {self.calibration_mode}
- **标定时间**: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}
- **标定数据对**: {len(self.calibrator.calibration_data)}

## 标定板参数
- **标定板尺寸**: {self.calibrator.board_width}mm × {self.calibrator.board_height}mm
- **圆形数量**: {len(self.calibrator.object_points)}个
- **圆形直径**: {self.calibrator.circle_diameter}mm

## 标定结果
"""
        
        if self.calibrator.hand_eye_transform is not None:
            report += f"""### 变换矩阵
```python
import numpy as np

# 手眼变换矩阵 ({self.calibration_mode})
hand_eye_transform = np.array({self.calibrator.hand_eye_transform.tolist()})
```

### 变换矩阵数值
{self.calibrator.hand_eye_transform}
"""
        
        # 添加验证结果
        validation = self.calibrator.validate_calibration()
        if 'error' not in validation:
            report += f"""
### 验证结果
- **平均误差**: {validation['mean_error']:.3f}m
- **标准差**: {validation['std_error']:.3f}m
- **最大误差**: {validation['max_error']:.3f}m
- **最小误差**: {validation['min_error']:.3f}m
- **中位数误差**: {validation['median_error']:.3f}m
- **样本数量**: {validation['num_samples']}

### 精度评估
"""
            if validation['mean_error'] < 0.005:  # 5mm
                report += "- **精度等级**: 优秀 (<5mm)\n"
            elif validation['mean_error'] < 0.01:  # 10mm
                report += "- **精度等级**: 良好 (5-10mm)\n"
            else:
                report += "- **精度等级**: 一般 (>10mm)\n"
        
        report += f"""
## 使用说明

### Eye-in-Hand模式 (AX=ZB)
- 相机安装在机械臂末端
- 变换矩阵将相机坐标转换为机械臂末端坐标
- 使用方法: `robot_point = hand_eye_transform @ camera_point_homogeneous`

### Eye-to-Hand模式 (AX=XB)
- 相机固定，机械臂移动
- 变换矩阵将相机坐标转换为机械臂基座坐标
- 使用方法: `robot_point = hand_eye_transform @ camera_point_homogeneous`

## 标定数据详情
"""
        
        for i, data in enumerate(self.calibrator.calibration_data):
            report += f"""
### 标定点 {i+1}
- **图像**: {os.path.basename(data['image_path'])}
- **机械臂位姿**: {data['robot_pose']}
- **时间戳**: {data['timestamp']}
"""
        
        with open(output_path, 'w', encoding='utf-8') as f:
            f.write(report)
        
        print(f"📄 标定报告已保存: {output_path}")

def main():
    """主函数"""
    # 用户提供的图像路径
    image_folder = r"C:\Users\Administrator\Desktop\相机图片标定板"
    
    # 如果Windows路径不可用，尝试Linux路径
    if not os.path.exists(image_folder):
        image_folder = "/mnt/c/Users/Administrator/Desktop/相机图片标定板"
    
    print(f"🚀 开始EasyHandEye标定 (使用现有图像)")
    print(f"📁 图像文件夹: {image_folder}")
    
    # 创建标定器 (Eye-in-Hand模式)
    calibrator = ExistingImagesCalibrator(calibration_mode='AX=ZB')
    
    try:
        # 执行标定
        success = calibrator.calibrate_with_existing_images(image_folder)
        
        if success:
            print(f"\n🎉 标定完成!")
            
            # 保存标定报告
            calibrator.save_calibration_report()
            
            print(f"\n📁 结果文件位置:")
            print(f"   - 变换矩阵: {os.path.join(calibrator.calibrator.output_dir, 'hand_eye_transform.npy')}")
            print(f"   - 标定结果: {os.path.join(calibrator.calibrator.output_dir, 'calibration_results.json')}")
            print(f"   - 标定报告: {os.path.join(calibrator.calibrator.output_dir, 'calibration_report.md')}")
            
        else:
            print(f"\n❌ 标定失败")
            
    except Exception as e:
        print(f"❌ 标定过程出错: {e}")
        import traceback
        traceback.print_exc()

if __name__ == "__main__":
    main()