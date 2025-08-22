#!/usr/bin/env python3
"""
简化的Eye-in-Hand手眼标定 - 纯平移版本
专门用于只需要平移变换的应用场景
忽略旋转，只计算相机坐标系到工具坐标系的平移偏移
"""

import numpy as np
from typing import List, Tuple
import matplotlib.pyplot as plt

class SimpleTranslationCalibration:
    def __init__(self):
        """初始化简化的手眼标定"""
        self.name = "Eye-in-Hand纯平移标定"
        
    def calculate_translation_offset(self, camera_points: List[Tuple], tcp_points: List[Tuple]) -> Tuple[np.ndarray, dict]:
        """
        计算相机坐标系到TCP坐标系的纯平移偏移
        
        Args:
            camera_points: 相机坐标系中的点列表 [(x, y, z), ...]，单位mm
            tcp_points: 对应的TCP坐标系中的点列表 [(x, y, z), ...]，单位mm
            
        Returns:
            (平移向量, 统计信息)
        """
        if len(camera_points) != len(tcp_points):
            raise ValueError("相机点和TCP点数量必须相同")
        
        if len(camera_points) < 3:
            raise ValueError("至少需要3个对应点")
        
        print(f"🎯 {self.name}")
        print("=" * 60)
        print(f"使用{len(camera_points)}个对应点计算平移偏移")
        
        # 转换为numpy数组
        camera_array = np.array(camera_points)
        tcp_array = np.array(tcp_points)
        
        print(f"\n📊 输入数据分析:")
        print(f"相机坐标范围:")
        print(f"  X: {camera_array[:, 0].min():.1f} ~ {camera_array[:, 0].max():.1f} mm")
        print(f"  Y: {camera_array[:, 1].min():.1f} ~ {camera_array[:, 1].max():.1f} mm") 
        print(f"  Z: {camera_array[:, 2].min():.1f} ~ {camera_array[:, 2].max():.1f} mm")
        
        print(f"\nTCP坐标范围:")
        print(f"  X: {tcp_array[:, 0].min():.1f} ~ {tcp_array[:, 0].max():.1f} mm")
        print(f"  Y: {tcp_array[:, 1].min():.1f} ~ {tcp_array[:, 1].max():.1f} mm")
        print(f"  Z: {tcp_array[:, 2].min():.1f} ~ {tcp_array[:, 2].max():.1f} mm")
        
        # 方法1：简单平均法
        print(f"\n🔧 方法1：简单平均偏移")
        differences = tcp_array - camera_array
        translation_avg = np.mean(differences, axis=0)
        
        print(f"各点的偏移量:")
        for i, diff in enumerate(differences):
            print(f"  点{i+1}: ({diff[0]:7.1f}, {diff[1]:7.1f}, {diff[2]:7.1f}) mm")
        
        print(f"平均偏移: ({translation_avg[0]:7.1f}, {translation_avg[1]:7.1f}, {translation_avg[2]:7.1f}) mm")
        
        # 方法2：最小二乘法（对于纯平移也就是平均值）
        print(f"\n🔧 方法2：最小二乘拟合")
        # 对于纯平移变换，最小二乘解就是平均值
        translation_lsq = np.mean(differences, axis=0)
        print(f"最小二乘偏移: ({translation_lsq[0]:7.1f}, {translation_lsq[1]:7.1f}, {translation_lsq[2]:7.1f}) mm")
        
        # 误差分析
        print(f"\n📊 误差分析:")
        errors = []
        for i in range(len(camera_points)):
            predicted_tcp = camera_array[i] + translation_avg
            actual_tcp = tcp_array[i]
            error = np.linalg.norm(predicted_tcp - actual_tcp)
            errors.append(error)
            print(f"  点{i+1} 误差: {error:.1f} mm")
        
        avg_error = np.mean(errors)
        max_error = np.max(errors)
        min_error = np.min(errors)
        std_error = np.std(errors)
        
        print(f"\n误差统计:")
        print(f"  平均误差: {avg_error:.1f} mm")
        print(f"  最大误差: {max_error:.1f} mm")
        print(f"  最小误差: {min_error:.1f} mm")
        print(f"  标准差: {std_error:.1f} mm")
        
        # 评估标定质量
        print(f"\n🎯 标定质量评估:")
        if avg_error < 20:
            print(f"  ✅ 优秀 (平均误差 < 20mm)")
        elif avg_error < 50:
            print(f"  ✅ 良好 (平均误差 < 50mm)")
        elif avg_error < 100:
            print(f"  ⚠️ 可接受 (平均误差 < 100mm)")
        else:
            print(f"  ❌ 需要改进 (平均误差 > 100mm)")
        
        # 构建变换矩阵（仅平移）
        T_cam2tcp = np.eye(4)
        T_cam2tcp[:3, 3] = translation_avg
        
        print(f"\n🎯 最终结果:")
        print(f"相机到TCP的平移偏移: ({translation_avg[0]:7.1f}, {translation_avg[1]:7.1f}, {translation_avg[2]:7.1f}) mm")
        print(f"变换矩阵（仅平移）:")
        print(T_cam2tcp)
        
        print(f"\n💡 使用方法:")
        print(f"tcp_point = camera_point + translation_offset")
        print(f"或者使用齐次坐标: tcp_point = T_cam2tcp @ camera_point_homogeneous")
        
        # 返回结果
        stats = {
            'translation_offset': translation_avg,
            'transform_matrix': T_cam2tcp,
            'avg_error': avg_error,
            'max_error': max_error,
            'min_error': min_error,
            'std_error': std_error,
            'errors': errors,
            'num_points': len(camera_points)
        }
        
        return translation_avg, stats
    
    def validate_calibration(self, translation_offset: np.ndarray, camera_points: List[Tuple], tcp_points: List[Tuple]):
        """验证标定结果"""
        print(f"\n🔍 标定结果验证:")
        print("-" * 40)
        
        for i, (cam_pt, tcp_pt) in enumerate(zip(camera_points, tcp_points)):
            predicted_tcp = np.array(cam_pt) + translation_offset
            actual_tcp = np.array(tcp_pt)
            error = np.linalg.norm(predicted_tcp - actual_tcp)
            
            print(f"验证点{i+1}:")
            print(f"  相机坐标: ({cam_pt[0]:7.1f}, {cam_pt[1]:7.1f}, {cam_pt[2]:7.1f})")
            print(f"  预测TCP:  ({predicted_tcp[0]:7.1f}, {predicted_tcp[1]:7.1f}, {predicted_tcp[2]:7.1f})")
            print(f"  实际TCP:  ({actual_tcp[0]:7.1f}, {actual_tcp[1]:7.1f}, {actual_tcp[2]:7.1f})")
            print(f"  误差: {error:.1f} mm {'✅' if error < 50 else '⚠️'}")
            print()

def main():
    """主函数：使用现有手动标定点进行简化标定"""
    
    # 使用quick_pixel_query.py中的手动标定点
    manual_calibration_data = [
        # 格式: (相机坐标mm, TCP坐标mm)
        ((58.8, 48.9, 247.0), (-290.9, 32.3, -393.5)),    # num:1
        ((81.9, 43.1, 353.0), (-282.9, 34.2, -486.1)),    # num:2  
        ((46.8, 119.0, 344.0), (-243.4, 78.5, -472.3)),   # num:3
        ((76.7, 88.5, 295.0), (-255.0, 159.1, -441.1)),   # num:4
        ((97.7, 85.0, 373.0), (-255.1, -41.3, -498.3)),   # num:5
        ((-53.0, 95.5, 327.0), (-255.4, 135.5, -437.0)),  # num:6
        ((-55.5, 101.7, 391.0), (-252.4, 157.7, -506.3)), # num:7
        ((35.7, 90.5, 397.0), (-252.4, 44.1, -516.9)),    # num:8
        ((241.8, 70.1, 403.0), (-243.4, -203.0, -532.2)), # num:9
        ((148.7, 80.6, 448.0), (-248.5, -73.6, -560.1))   # num:10
    ]
    
    # 分离相机点和TCP点
    camera_points = [data[0] for data in manual_calibration_data]
    tcp_points = [data[1] for data in manual_calibration_data]
    
    # 创建标定器
    calibrator = SimpleTranslationCalibration()
    
    # 执行简化标定
    translation_offset, stats = calibrator.calculate_translation_offset(camera_points, tcp_points)
    
    # 验证结果
    calibrator.validate_calibration(translation_offset, camera_points, tcp_points)
    
    # 与现有变换矩阵对比
    print(f"\n📊 与现有复杂变换矩阵对比:")
    print("-" * 60)
    
    # 现有变换矩阵
    current_transform = np.array([
        [-0.233311,  -0.865085,   0.444064,     -329.8],
        [-0.972278,   0.200238,  -0.120748,      125.2],
        [ 0.015539,  -0.459926,  -0.887821,     -129.9],
        [       0.0,        0.0,        0.0,        1.0]
    ])
    
    # 比较精度
    current_errors = []
    simple_errors = []
    
    for cam_pt, tcp_pt in zip(camera_points, tcp_points):
        # 现有变换矩阵预测
        cam_homo = np.array([cam_pt[0], cam_pt[1], cam_pt[2], 1])
        current_pred = current_transform @ cam_homo
        current_error = np.linalg.norm(current_pred[:3] - np.array(tcp_pt))
        current_errors.append(current_error)
        
        # 简化变换预测
        simple_pred = np.array(cam_pt) + translation_offset
        simple_error = np.linalg.norm(simple_pred - np.array(tcp_pt))
        simple_errors.append(simple_error)
    
    print(f"现有复杂变换矩阵:")
    print(f"  平均误差: {np.mean(current_errors):.1f} mm")
    print(f"  最大误差: {np.max(current_errors):.1f} mm")
    
    print(f"\n简化纯平移变换:")
    print(f"  平均误差: {np.mean(simple_errors):.1f} mm")
    print(f"  最大误差: {np.max(simple_errors):.1f} mm")
    
    if np.mean(simple_errors) < np.mean(current_errors):
        print(f"  ✅ 简化方法精度更高！")
    else:
        print(f"  ⚠️ 复杂方法精度更高")
    
    # 保存结果
    print(f"\n💾 保存简化标定结果:")
    
    # 保存numpy格式
    np.save('simple_translation_offset.npy', translation_offset)
    
    # 保存文本格式
    with open('simple_calibration_result.txt', 'w', encoding='utf-8') as f:
        f.write("Eye-in-Hand 简化纯平移标定结果\n")
        f.write("=" * 50 + "\n\n")
        
        f.write("标定方法: 纯平移偏移计算\n")
        f.write("应用场景: 机械臂只做平移运动，不改变姿态\n\n")
        
        f.write(f"相机到TCP的平移偏移 (单位: mm):\n")
        f.write(f"X偏移: {translation_offset[0]:8.1f} mm\n")
        f.write(f"Y偏移: {translation_offset[1]:8.1f} mm\n")
        f.write(f"Z偏移: {translation_offset[2]:8.1f} mm\n\n")
        
        f.write(f"标定精度:\n")
        f.write(f"平均误差: {stats['avg_error']:.1f} mm\n")
        f.write(f"最大误差: {stats['max_error']:.1f} mm\n")
        f.write(f"标准差: {stats['std_error']:.1f} mm\n\n")
        
        f.write("Python代码使用示例:\n")
        f.write("import numpy as np\n\n")
        f.write("# 简化的平移偏移\n")
        f.write(f"translation_offset = np.array([{translation_offset[0]:.1f}, {translation_offset[1]:.1f}, {translation_offset[2]:.1f}])\n\n")
        f.write("# 使用方法\n")
        f.write("# tcp_point = camera_point + translation_offset\n")
        f.write("# 例如: tcp_pos = np.array([cam_x, cam_y, cam_z]) + translation_offset\n")
    
    print(f"  ✅ 平移偏移向量: simple_translation_offset.npy")
    print(f"  ✅ 标定结果摘要: simple_calibration_result.txt")
    
    print(f"\n🎯 最终推荐:")
    print(f"平移偏移: ({translation_offset[0]:7.1f}, {translation_offset[1]:7.1f}, {translation_offset[2]:7.1f}) mm")
    print(f"平均精度: {stats['avg_error']:.1f} mm")
    print(f"适用于: 机械臂纯平移运动的抓取任务")

if __name__ == "__main__":
    main()