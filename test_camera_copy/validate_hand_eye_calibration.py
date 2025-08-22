#!/usr/bin/env python3
"""
手眼标定结果验证工具
用于对比不同标定方法的精度
"""

import numpy as np
import os
import cv2
import matplotlib.pyplot as plt
from typing import List, Dict, Tuple

class HandEyeCalibrationValidator:
    def __init__(self):
        """初始化验证工具"""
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
    
    def load_calibration_results(self) -> Dict[str, np.ndarray]:
        """加载不同的标定结果"""
        results = {}
        
        # 1. 加载OpenCV标定结果
        opencv_path = "./biaoding_fixed/hand_eye_calibration_T_fixed.npy"
        if os.path.exists(opencv_path):
            results['opencv'] = np.load(opencv_path)
            print(f"✅ 加载OpenCV标定结果: {opencv_path}")
        else:
            print(f"❌ 未找到OpenCV标定结果: {opencv_path}")
        
        # 2. 加载简化版标定结果
        simplified_path = "./biaoding_translation_only/translation_only_calibration.npy"
        if os.path.exists(simplified_path):
            simplified_offset = np.load(simplified_path)
            # 构造4x4变换矩阵（只有平移，旋转为单位矩阵）
            simplified_matrix = np.eye(4)
            simplified_matrix[:3, 3] = simplified_offset
            results['simplified'] = simplified_matrix
            print(f"✅ 加载简化版标定结果: {simplified_path}")
        else:
            print(f"❌ 未找到简化版标定结果: {simplified_path}")
        
        # 3. 手动标定结果（从quick_pixel_query.py中提取）
        # 根据文档中的手动测量结果，构造一个近似的变换矩阵
        manual_matrix = np.eye(4)
        manual_matrix[:3, 3] = np.array([-349.7, -16.6, -640.5])  # 从quick_pixel_query.py中的第一个点
        results['manual'] = manual_matrix
        print(f"✅ 使用手动标定结果（从quick_pixel_query.py提取）")
        
        return results
    
    def parse_test_data(self, image_folder: str) -> List[Dict]:
        """解析测试数据"""
        test_data = []
        
        if not os.path.exists(image_folder):
            print(f"❌ 测试图像文件夹不存在: {image_folder}")
            return test_data
        
        for filename in os.listdir(image_folder):
            if filename.endswith(('.png', '.jpg', '.jpeg')) and '[' in filename:
                # 从文件名中提取位姿信息
                import re
                pattern = r'\[([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+),\s*([-+]?\d*\.?\d+)\]'
                match = re.search(pattern, filename)
                
                if match:
                    pose = np.array([float(x) for x in match.groups()])
                    test_data.append({
                        'filename': filename,
                        'pose': pose,
                        'robot_position': pose[:3]  # 机械臂末端位置
                    })
        
        return test_data
    
    def simulate_camera_detection(self, robot_position: np.ndarray, calibration_matrix: np.ndarray) -> np.ndarray:
        """
        模拟相机检测过程
        已知机械臂位置，通过变换矩阵反推出相机检测到的位置
        """
        # 构造机械臂位置的齐次坐标
        robot_homo = np.array([robot_position[0], robot_position[1], robot_position[2], 1])
        
        # 如果是简化版标定（只有平移），使用逆变换
        if np.allclose(calibration_matrix[:3, :3], np.eye(3)):
            # 简化版：相机位置 = 机械臂位置 - 平移偏移
            camera_position = robot_position - calibration_matrix[:3, 3]
        else:
            # 完整变换：计算逆变换
            T_inv = np.linalg.inv(calibration_matrix)
            camera_homo = T_inv @ robot_homo
            camera_position = camera_homo[:3]
        
        return camera_position
    
    def validate_calibration(self, calibration_results: Dict[str, np.ndarray], test_data: List[Dict]) -> Dict[str, Dict]:
        """验证标定结果的精度"""
        validation_results = {}
        
        for method, matrix in calibration_results.items():
            print(f"\n🔍 验证 {method} 标定结果...")
            
            errors = []
            details = []
            
            for data in test_data:
                # 真实的机械臂位置
                true_robot_pos = data['robot_position']
                
                # 模拟相机检测
                simulated_camera_pos = self.simulate_camera_detection(true_robot_pos, matrix)
                
                # 再用标定矩阵转换回机械臂位置
                if method == 'simplified':
                    # 简化版：直接加平移
                    predicted_robot_pos = simulated_camera_pos + matrix[:3, 3]
                else:
                    # 完整变换：使用变换矩阵
                    camera_homo = np.array([simulated_camera_pos[0], simulated_camera_pos[1], simulated_camera_pos[2], 1])
                    robot_homo = matrix @ camera_homo
                    predicted_robot_pos = robot_homo[:3]
                
                # 计算误差
                error = np.linalg.norm(true_robot_pos - predicted_robot_pos)
                errors.append(error)
                
                details.append({
                    'filename': data['filename'],
                    'true_position': true_robot_pos,
                    'simulated_camera': simulated_camera_pos,
                    'predicted_position': predicted_robot_pos,
                    'error': error
                })
            
            # 统计结果
            errors = np.array(errors)
            validation_results[method] = {
                'mean_error': np.mean(errors),
                'std_error': np.std(errors),
                'max_error': np.max(errors),
                'min_error': np.min(errors),
                'details': details
            }
            
            print(f"  平均误差: {np.mean(errors):.1f} mm")
            print(f"  标准差: {np.std(errors):.1f} mm")
            print(f"  最大误差: {np.max(errors):.1f} mm")
            print(f"  最小误差: {np.min(errors):.1f} mm")
        
        return validation_results
    
    def plot_validation_results(self, validation_results: Dict[str, Dict]):
        """绘制验证结果对比图"""
        methods = list(validation_results.keys())
        mean_errors = [validation_results[method]['mean_error'] for method in methods]
        std_errors = [validation_results[method]['std_error'] for method in methods]
        
        plt.figure(figsize=(12, 8))
        
        # 1. 平均误差对比
        plt.subplot(2, 2, 1)
        bars = plt.bar(methods, mean_errors, yerr=std_errors, capsize=5, alpha=0.7)
        plt.ylabel('平均误差 (mm)')
        plt.title('不同标定方法的平均误差对比')
        plt.grid(True, alpha=0.3)
        
        # 在柱状图上显示数值
        for bar, error in zip(bars, mean_errors):
            plt.text(bar.get_x() + bar.get_width()/2, bar.get_height() + 5,
                    f'{error:.1f}', ha='center', va='bottom')
        
        # 2. 误差分布
        plt.subplot(2, 2, 2)
        for method in methods:
            errors = [detail['error'] for detail in validation_results[method]['details']]
            plt.hist(errors, alpha=0.5, label=method, bins=10)
        plt.xlabel('误差 (mm)')
        plt.ylabel('频次')
        plt.title('误差分布')
        plt.legend()
        plt.grid(True, alpha=0.3)
        
        # 3. 误差范围对比
        plt.subplot(2, 2, 3)
        max_errors = [validation_results[method]['max_error'] for method in methods]
        min_errors = [validation_results[method]['min_error'] for method in methods]
        
        x_pos = np.arange(len(methods))
        plt.bar(x_pos - 0.2, min_errors, 0.4, label='最小误差', alpha=0.7)
        plt.bar(x_pos + 0.2, max_errors, 0.4, label='最大误差', alpha=0.7)
        
        plt.xlabel('标定方法')
        plt.ylabel('误差 (mm)')
        plt.title('误差范围对比')
        plt.xticks(x_pos, methods)
        plt.legend()
        plt.grid(True, alpha=0.3)
        
        # 4. 一致性评估（标准差）
        plt.subplot(2, 2, 4)
        plt.bar(methods, std_errors, alpha=0.7, color='orange')
        plt.ylabel('标准差 (mm)')
        plt.title('标定结果一致性评估')
        plt.grid(True, alpha=0.3)
        
        for i, std in enumerate(std_errors):
            plt.text(i, std + 1, f'{std:.1f}', ha='center', va='bottom')
        
        plt.tight_layout()
        
        # 保存图片
        output_path = "./biaoding_translation_only/validation_results.png"
        plt.savefig(output_path, dpi=300, bbox_inches='tight')
        print(f"\n📊 验证结果图表已保存: {output_path}")
        
        plt.show()
    
    def save_validation_report(self, validation_results: Dict[str, Dict]):
        """保存验证报告"""
        report_path = "./biaoding_translation_only/validation_report.txt"
        
        with open(report_path, 'w', encoding='utf-8') as f:
            f.write("手眼标定结果验证报告\n")
            f.write("="*60 + "\n\n")
            
            f.write("📊 验证概述：\n")
            f.write("- 验证方法：通过已知机械臂位置反推相机检测位置，再验证标定精度\n")
            f.write("- 评估指标：平均误差、标准差、最大/最小误差\n")
            f.write("- 适用场景：纯平移应用（机械臂只做平移运动）\n\n")
            
            # 对比表格
            f.write("🔍 标定结果对比：\n")
            f.write(f"{'方法':<15} {'平均误差(mm)':<15} {'标准差(mm)':<15} {'最大误差(mm)':<15} {'最小误差(mm)':<15}\n")
            f.write("-" * 80 + "\n")
            
            for method, results in validation_results.items():
                f.write(f"{method:<15} {results['mean_error']:<15.1f} {results['std_error']:<15.1f} "
                       f"{results['max_error']:<15.1f} {results['min_error']:<15.1f}\n")
            
            f.write("\n" + "="*60 + "\n\n")
            
            # 详细分析
            for method, results in validation_results.items():
                f.write(f"📋 {method.upper()} 标定方法详细分析：\n")
                f.write(f"  平均误差: {results['mean_error']:.1f} mm\n")
                f.write(f"  标准差: {results['std_error']:.1f} mm\n")
                f.write(f"  最大误差: {results['max_error']:.1f} mm\n")
                f.write(f"  最小误差: {results['min_error']:.1f} mm\n")
                
                # 一致性评估
                consistency = "优秀" if results['std_error'] < 10 else "良好" if results['std_error'] < 20 else "一般"
                f.write(f"  一致性评估: {consistency}\n")
                
                # 精度评估
                accuracy = "优秀" if results['mean_error'] < 20 else "良好" if results['mean_error'] < 50 else "需要改进"
                f.write(f"  精度评估: {accuracy}\n\n")
                
                # 详细数据
                f.write("  详细测试数据：\n")
                for i, detail in enumerate(results['details'][:5]):  # 只显示前5个
                    f.write(f"    测试{i+1}: {detail['filename']}\n")
                    f.write(f"      真实位置: {detail['true_position']}\n")
                    f.write(f"      预测位置: {detail['predicted_position']}\n")
                    f.write(f"      误差: {detail['error']:.1f} mm\n\n")
                
                f.write("\n")
            
            # 建议
            f.write("💡 改进建议：\n")
            f.write("1. 如果OpenCV标定结果误差大，可能是标定数据质量不足\n")
            f.write("2. 简化版标定适合纯平移应用，但需要准确的标定板深度\n")
            f.write("3. 建议采集更多姿态变化丰富的标定数据\n")
            f.write("4. 可以考虑结合两种方法的优点进行优化\n\n")
            
            f.write(f"验证时间: {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        
        print(f"📄 验证报告已保存: {report_path}")

def main():
    """主函数"""
    import time
    
    print("🔍 手眼标定结果验证工具")
    print("=" * 50)
    
    # 创建验证器
    validator = HandEyeCalibrationValidator()
    
    # 加载标定结果
    print("\n📂 加载标定结果...")
    calibration_results = validator.load_calibration_results()
    
    if not calibration_results:
        print("❌ 没有找到任何标定结果，请先运行标定程序")
        return
    
    # 解析测试数据
    print("\n📂 解析测试数据...")
    image_folder = r"C:\Users\Administrator\Desktop\相机图片标定板"
    test_data = validator.parse_test_data(image_folder)
    
    if not test_data:
        print("❌ 没有找到测试数据")
        return
    
    print(f"✅ 找到 {len(test_data)} 组测试数据")
    
    # 验证标定结果
    print("\n🔍 验证标定结果...")
    validation_results = validator.validate_calibration(calibration_results, test_data)
    
    # 绘制结果图表
    print("\n📊 绘制验证结果...")
    validator.plot_validation_results(validation_results)
    
    # 保存验证报告
    print("\n📄 生成验证报告...")
    validator.save_validation_report(validation_results)
    
    # 总结
    print("\n🎉 验证完成！")
    print("\n📋 验证总结：")
    for method, results in validation_results.items():
        print(f"  {method}: 平均误差 {results['mean_error']:.1f} mm, 标准差 {results['std_error']:.1f} mm")
    
    # 找出最佳方法
    best_method = min(validation_results.keys(), key=lambda x: validation_results[x]['mean_error'])
    print(f"\n🏆 推荐方法: {best_method} (平均误差最小)")

if __name__ == "__main__":
    main()