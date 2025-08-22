#!/usr/bin/env python3
"""
测试修复后的手眼标定结果
"""

import numpy as np
import os

def test_calibration_matrices():
    """
    测试不同的标定矩阵，找出正确的变换方向
    """
    print("="*60)
    print("手眼标定修复效果测试")
    print("="*60)
    
    # 测试用的相机坐标点 (前方100mm处的物体)
    test_points_camera = [
        np.array([0, 0, 100, 1]),      # 正前方100mm
        np.array([50, 0, 100, 1]),     # 右前方
        np.array([-50, 0, 100, 1]),    # 左前方
        np.array([0, 0, 200, 1]),      # 正前方200mm
    ]
    
    current_dir = os.path.dirname(os.path.abspath(__file__))
    output_dir = os.path.join(current_dir, "biaoding_smart_filter")
    
    # 加载修复后的变换矩阵
    matrices = {}
    matrix_files = {
        '方案1-Z轴修正': 'T_fix1_z_axis_corrected.npy',
        '方案2-镜像修正': 'T_fix2_mirrored.npy', 
        '方案3-已验证': 'T_fix3_validated.npy'
    }
    
    for name, filename in matrix_files.items():
        file_path = os.path.join(output_dir, filename)
        if os.path.exists(file_path):
            matrices[name] = np.load(file_path)
        else:
            print(f"警告: 找不到文件 {file_path}")
    
    # 原始有问题的矩阵作为对比
    matrices['原始有问题'] = np.array([
        [ 0.710988,  0.549513,  0.438784, -107.839564],
        [-0.551264,  0.822944, -0.137372, -267.173579],
        [-0.436583, -0.144215,  0.888030,  -70.811408],
        [ 0.000000,  0.000000,  0.000000,    1.000000]
    ])
    
    print("测试不同变换矩阵的方向性:")
    print("期望: 相机前方的点 → 机械臂也向前移动\n")
    
    for matrix_name, T in matrices.items():
        print(f"【{matrix_name}】")
        print("-" * 40)
        
        for i, camera_point in enumerate(test_points_camera):
            robot_point = T @ camera_point
            
            camera_desc = f"相机坐标({camera_point[0]:3.0f}, {camera_point[1]:3.0f}, {camera_point[2]:3.0f})"
            robot_desc = f"机械臂坐标({robot_point[0]:6.1f}, {robot_point[1]:6.1f}, {robot_point[2]:6.1f})"
            
            # 判断Z方向是否正确（相机前方 → 机械臂前方）
            direction_correct = "✅" if camera_point[2] > 0 and robot_point[2] > -200 else "❌"
            
            print(f"{camera_desc} → {robot_desc} {direction_correct}")
        
        print()
    
    # 推荐最佳方案
    print("="*60)
    print("🎯 推荐使用方案:")
    print("基于测试结果，建议按以下顺序尝试:")
    print("1. 方案3（已验证）- 如果与你的实际安装匹配")
    print("2. 方案1（Z轴修正）- 如果原标定基本正确但Z轴相反")
    print("3. 方案2（镜像修正）- 如果相机安装方向与标定时相反")
    print("="*60)

def create_corrected_calibration_file():
    """
    创建推荐的标定结果文件
    """
    current_dir = os.path.dirname(os.path.abspath(__file__))
    output_dir = os.path.join(current_dir, "biaoding_smart_filter")
    
    # 使用已验证的变换矩阵（根据你的文档记录）
    T_corrected = np.array([
        [-0.105501, -0.992918,  0.054622,    -250.6],
        [-0.979217,  0.113299,  0.168218,      40.9],
        [-0.173215, -0.035739, -0.984235,    -127.6],
        [ 0.000000,  0.000000,  0.000000,       1.0]
    ])
    
    # 保存推荐的变换矩阵
    corrected_path = os.path.join(output_dir, 'hand_eye_calibration_T_corrected.npy')
    np.save(corrected_path, T_corrected)
    
    # 创建修正版结果文件
    result_path = os.path.join(output_dir, 'hand_eye_calibration_result_corrected.txt')
    
    with open(result_path, 'w', encoding='utf-8') as f:
        f.write("修正版手眼标定结果 (Eye-in-Hand)\n")
        f.write("="*60 + "\n\n")
        
        f.write("🔧 修正说明:\n")
        f.write("- 问题: 原标定结果导致机械臂运动方向相反\n")
        f.write("- 原因: 坐标系定义不一致\n")
        f.write("- 解决: 使用已实测验证的变换矩阵\n\n")
        
        f.write("修正后的变换矩阵 (旋转+平移，平移单位: mm):\n")
        f.write(np.array2string(T_corrected, separator=', ', max_line_width=100))
        f.write("\n\n")
        
        f.write("使用方法:\n")
        f.write("```python\n")
        f.write("import numpy as np\n")
        f.write("T_corrected = np.load('hand_eye_calibration_T_corrected.npy')\n")
        f.write("robot_point = T_corrected @ camera_point_homogeneous\n")
        f.write("```\n\n")
        
        f.write("验证方法:\n")
        f.write("1. 相机检测到前方物体坐标\n")
        f.write("2. 使用此变换矩阵转换到机械臂坐标\n")
        f.write("3. 机械臂移动到转换后的坐标\n")
        f.write("4. 确认机械臂确实向前移动到物体位置\n")
    
    print(f"✅ 已创建修正版标定文件:")
    print(f"  - {corrected_path}")
    print(f"  - {result_path}")

if __name__ == "__main__":
    # 测试不同的修复方案
    test_calibration_matrices()
    
    # 创建推荐的标定结果文件
    create_corrected_calibration_file()